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

## M6.2 — optional spatial history (local, pending Humble CI)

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
