# M6.1 — optional acoustic metadata history

M6.1 implemented and software accepted on feat/m6-acoustic-memory
(8055e18, Humble CI 52481494995; 654 tests and real restart graph passed). Existing pipelines do not enable
recording by default. The memory consumer is independent of libaudition,
ODAS, speech models, Nav2 and PDDL; it consumes only canonical event metadata.

## Run after the normal audition pipeline

Use an owner-controlled private directory and a new database file.

```sh
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
mkdir -m 700 -p "$HOME/audition-history"
ros2 launch audition_bringup m6_memory.launch.py \
  database_path:="$HOME/audition-history/events.sqlite" \
  robot_id:=robot_a mode:=live clock_domain:=ros clock_epoch:=boot_001 \
  map_id:=office map_revision:=r1
ros2 service call /audition/memory/query_events audition_msgs/srv/QueryMemoryEvents \
  "{limit: 20, after_row_id: 0}"
ros2 service call /audition/memory/status audition_msgs/srv/GetMemoryStatus "{}"
```

Use `audition_namespace:=robot_a/audition` for a correspondingly
namespaced canonical scene. Select `mode:=replay` and a distinct explicit
clock epoch for each independent replay/time-reset run. With
`use_sim_time:=true`, specify `clock_domain:=simulation`. The clock
domain and epoch are operator-provided metadata, not inferred
synchronization. M6 remains history only. ROS clock rollback stops new admissions
until the operator restarts with a new epoch; changing map context requires
a restart. Runtime context changes are refused. No transform or metric
position is fabricated.

Records retain the original event and source identity, label/model/taxonomy,
score kind, interval and header stamp, latest transition, first/last wall
ingestion times, and the explicit robot/namespace/mode/clock/map context.
The event record is the latest accepted state (not an immutable log of
every UPDATE). A missing STARTED produces `started_seen=false`, not an
invented start. Crashes leave open events open. Canonical stream cursors
reject duplicated or reordered sequence numbers, even after retention.
Within retained history a terminal event cannot be restarted. Cursor
admission assumes the single canonical scene publisher owns its session and
sequence; a newly minted later-sequence fake transition is not authentic
historical evidence. ROS DDS is not an authentication boundary.

Query is exact-context only, optional class/session filter. Request page
size 1–100 and repeat using `next_after_row_id` until no records. Each page
is a bounded SQLite read snapshot; across pages concurrent retention or
updates can change the results. No arbitrary SQL, no transcript text,
audio, speaker biometrics or inferred metric location. Existing legacy
topics remain unchanged.

## Resource bounds and retention

Node startup defaults: queue 128, max rows 10,000, stream cursors 2,048,
age 30 days, budget 64 MiB. Override the node parameters directly when
needed. Old rows in the configured context are pruned by ingestion wall
time (periodic housekeeping); at row capacity the oldest terminal records
in that context are evicted, never marked ended by eviction. If only open
records remain, refuse new events rather than quietly dropping history.
Stream cursors remain to prevent replays, and exhaustion refuses new
sessions until an operator rotates the database. Database page growth is
limited to half the configured budget, leaving WAL space; actual DB/WAL/SHM
bytes are measured before new writes. SQLite/WAL can transiently exceed the
threshold during transactions or external reader activity: this is an
admission threshold, not a filesystem quota. Backpressure, capacity rejects,
write failures, duplicates and retention counts are visible in status.
No blocking database I/O in the subscription callback; SQLite queries run
on their own short-lived read connection. One writer joins on shutdown.
Use an owner-only database (new files are 0600). Only expose the query
service on a trusted ROS network. Storage/retention policy is operator
controlled; never interpret historical events as current presence.

## Verification

```sh
python3 -m unittest discover -s audition_memory/test -v
```

The actual Humble workflow also launches the existing C++ canonical
scene with deterministic injected source/event metadata, tests
DDS transport to the new memory node, queries the terminal event, restarts
the memory process and queries the same committed record. This does not
test model accuracy, real sound, HIL or a real-world robot.

## M6.2 — optional spatial history (Humble CI software PASS)

The node remains opt-in. To enable exact-time observer pose, configure
`observer_frame:=base_link map_frame:=map zones_path:=/absolute/zones.json`.
The ROS clock domain must match `use_sim_time`. Example zone config:

```json
{"map_id":"office","map_revision":"r1","frame":"map",
 "zones":[{"id":"kitchen","polygon":[[0,0],[4,0],[4,4],[0,4]]},
          {"id":"office","polygon":[[5,0],[10,0],[10,4],[5,4]]}]}
```

Observer position/orientation comes from exact-time TF2 at the canonical
event's original `observed_start`, not the latest transform or its
publication time. Wait up to 350 ms on an ordered bounded queue (128
default; startup-only node parameters `tf_wait_ms` and
`pending_tf_depth`). Missing/unusable/zero-time TF yields an unavailable
observer, and a later valid event transition can fill missing historical
evidence at the same exact stamp. First accepted evidence per kind is
immutable. Evidence and event rows are stored separately and removed
together on retention. Clock rollback is fail-closed (epoch_invalid in
status); restart with a distinct epoch. Polygon configuration is fixed
within a map context; different map revision is a new partition.

No metric producer is assumed. A deployment may explicitly configure
`bearing_provider` and/or `metric_provider` and publish
`audition_msgs/msg/MemorySpatialEvidence` on
`/audition/memory/spatial_evidence`. Default empty provider IDs disable
these inputs. Provider messages must be independently validated by the
operator; this name allow-list is not DDS authentication. The exact
robot/namespace/mode/clock/epoch/map/revision, canonical event/session/
source generation, and original start stamp must match an already
admitted event. Inputs before their event are refused; providers can retry
after admission. Bearing is a unit vector and origin in its original frame;
it never supplies a source point or zone. A metric source must be in the
configured map frame with finite symmetric PSD covariance; its 2-sigma
XY uncertainty disk must not touch a zone boundary or overlap other
places to be labeled in a room. Unknown, outside, ambiguous and unconfigured
remain distinct. No diagnostic M4 topics subscribe to this interface;
a test fixture is not a verified real localization provider.

```sh
ros2 service call /audition/memory/query_events audition_msgs/srv/QueryMemoryEvents   "{limit: 20, heard_in_zone: kitchen, source_in_zone: office}"
ros2 service call /audition/memory/place_summary audition_msgs/srv/GetMemoryPlaceSummary   "{class_label: Speech}"
```

Room counts count distinct retained event records with each evidence
kind, not repeated UPDATEs or measured exposure. Heard-in and
source-in are independent; the same event can be heard in kitchen and
localized in office. Unassigned totals include missing/outside/ambiguous
evidence, and are not absence of sound. No motion, Nav2 or PDDL facts
are generated by this node.

## M6.3 — bounded pattern query (Humble software PASS)

The new read-only `/audition/memory/patterns` service
(`audition_msgs/srv/GetMemoryPatterns`) compares two disjoint half-open
ranges in one explicit context and exact class/taxonomy/model. Choose
`location_kind: 255` for all retained events, or `0` (heard in the
specified zone via observer TF), or `2` (independently localized source
in the specified zone). Location is attributed at event start, not
continuous occupancy. A bearing is not a source zone.

For each range, `distinct_events` counts retained records overlapping
the range, not lifecycle messages. `observed_duration_ns` sums clipped
observed intervals (overlapping events can contribute simultaneous
event-time, so the sum may exceed elapsed time). Incomplete starts,
cancellations and open records remain visible but do not count as
completed starts. Completions are counted once, by their original
start within the supplied exposure intervals, not by end or ingestion
time. Evidence IDs refer to those completed starts in retained history,
up to 100 IDs per window, with exact counts and a truncation flag.

Exposure is optional, never inferred from elapsed time or the presence
of events. A caller may provide known observed intervals for each range
and the requested class/model/place with a nonempty `exposure_provider`
identifier. Overlaps are merged; intervals must lie inside their range.
It is caller-reported metadata, not authenticated capture coverage.
Only when both exposure durations are supplied, both windows have at
least the requested `min_events` completed starts, and current
known ingestion/retention/epoch conditions permit it, the query compares:

    observed_rate = completed_starts / exposure_hours
    rate_ratio = current_rate / baseline_rate

Ratio at least `ratio_threshold` yields `increase`; at most its
reciprocal yields `decrease`; otherwise `no_threshold_crossing`.
The returned threshold and minimum evidence are explicit, with
`uncertainty: not_estimated`. This is a configurable descriptive heuristic, not a statistical
confidence interval or proof of a fault, hazard, absence of sound or
current source presence. Unavailable exposure, insufficient counts,
incomplete observations, known dropped/pruned rows, invalid epoch or
concurrent changing ingestion suppress the ratio advisory. Historical
loss before process restart is not reconstructible from existing
metadata; the rates remain conditional on supplied exposure and
retained history, not a completeness guarantee.

Example using seconds expressed as nanoseconds in a replay epoch:

```sh
ros2 service call /audition/memory/patterns audition_msgs/srv/GetMemoryPatterns \
  "{robot_id: robot-a, instance: /audition, mode: replay, clock_domain: simulation, clock_epoch: e1, map_id: office, map_revision: r1, class_label: Speech, taxonomy_version: tax-v1, model_id: model-v1, location_kind: 255, baseline_start_ns: 0, baseline_end_ns: 10000000000, current_start_ns: 10000000000, current_end_ns: 20000000000, min_events: 3, ratio_threshold: 2.0}"
```

This example deliberately has no exposure and therefore reports
counts/durations and `unknown_exposure`, not an inferred change.
For an independently observed replay interval, add both
`baseline_exposure` and `current_exposure` arrays of
`{start_ns, end_ns}` and the explicit provider identifier.
Use trusted ROS networks only. Maximum 31 days and 64 exposure
intervals per window, 4096 matching records per query, 200 ms SQLite
progress budget. Narrow an oversized query; no silent truncation of
statistics. No schema migration, learned model, periodic publication,
persistent proposal, PlanSys2 fact or movement command is introduced.

## M6.4 — explicit historical revisit advisory

Opt in with `revisit_enabled:=true` on the memory launch. This is a
read-only **advisory**, not a current source, validated navigation
destination, behavior trigger, motion permission, or PDDL fact. It is
available only with a matching authoritative ROS/simulation clock; the
context, frame, map revision, provider and epoch are startup configuration.

Use evidence row IDs from a retained-event query or M6.3 pattern result.
The caller selects the exact label/taxonomy/model and either OBSERVER
(0, the observed robot pose) or SOURCE (2, the separately verified
metric observation). The server looks them up in the configured context,
never uses the caller's coordinates or bearing-only diagnostics. All
IDs must still be retained in the same context and exact label/model.
Only complete STARTED→ENDED records with valid exact-start spatial
evidence, no future stamps, and within the requested bounded lookback
(1 ns–31 days) can contribute. SOURCE must match the configured metric
provider; a configured-provider name is not authentication. Ambiguous
and outside mapped locations are excluded. A known zone is deduplicated
within its kind; if polygons are unconfigured, only exactly identical
stored map-frame positions deduplicate. Rank by distinct selected
evidence count then most recent observed start; choose the latest actual
stored location, not a fabricated centroid. Counts describe selected
records only, not observation exposure, a recurrence estimate or a
statistical confidence. Incomplete, stale, missing or invalid spatial
evidence cannot count.

```sh
ros2 service call /audition/memory/revisit_proposals audition_msgs/srv/GetMemoryRevisitProposals \
  '{robot_id: robot, instance: /audition, mode: replay, clock_domain: simulation,
    clock_epoch: e1, map_id: office, map_revision: r1,
    class_label: Speech, taxonomy_version: fixture, model_id: fixture,
    location_kind: 0, evidence_ids: [1], lookback_ns: 20000000000,
    ttl_ms: 5000, max_proposals: 4}'
```

Replace evidence IDs and scope with real values from the same node. The
response contains its map context, observed timestamp and actual
`MemoryLocation`, reason, retained evidence IDs and expiry. Limits are
100 input evidence IDs, 16 proposals per query, 64 pending per node
(oldest evicted), with TTL 1–60000 ms. A proposal expires when either
the context clock or the server-local steady clock reaches the deadline;
pausing simulation cannot keep it alive indefinitely. Read-only selection
and acceptance recheck clocks after the DB query. The cache is ephemeral
and a restart, clock rollback, expired/pruned evidence, wrong context or
already-consumed ID cannot accept the earlier proposal.

An operator/client may explicitly acknowledge a returned proposal:

```sh
ros2 service call /audition/memory/accept_revisit audition_msgs/srv/AcceptMemoryRevisitProposal \
  '{robot_id: robot, instance: /audition, mode: replay, clock_domain: simulation,
    clock_epoch: e1, map_id: office, map_revision: r1,
    proposal_id: "<returned ID>"}'
```

Acceptance revalidates the retained evidence and returns the same proposal
once. An accepted proposal is still historical advice; it does not
publish a target, set a PDDL predicate, invoke Nav2, or authenticate a
caller. External navigation must verify current map/obstacles/reachability,
operator permissions and physical safety independently. The fixture is
replay metadata, not field-localization evidence. M6.4 native SQLite
tests pass; actual ROS graph acceptance pending CI.
