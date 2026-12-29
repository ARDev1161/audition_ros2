# M6.1 — optional acoustic metadata history

Implemented on feat/m6-acoustic-memory, software acceptance pending the
real Humble graph test and full CI. Existing pipelines do not enable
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
synchronization. M6.1 is history only; automatic clock-reset and map
change handling for live spatial caches belongs to M6.2. Restart the
memory consumer when changing context. Runtime changes to these parameters
are refused. No transform or metric/source position is fabricated.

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
