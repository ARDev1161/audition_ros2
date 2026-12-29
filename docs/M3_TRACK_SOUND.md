# M3 TrackSound — bounded advisory tracking

The optional `m3_track_sound.launch.py` starts a standalone `TrackSound` ROS 2
action server. It subscribes to namespaced `attention/target_base` from the
existing timestamped TF2 bridge and publishes **feedback only** for each
new valid observation during a bounded goal window. It never issues robot
motion, camera commands, Nav2 goals, or costmap changes.

```bash
ros2 launch audition_bringup m3_track_sound.launch.py audition_namespace:=robot_a/audition
ros2 action send_goal /robot_a/audition/track_sound audition_msgs/action/TrackSound \
  '{source_id: "", timeout_ms: 5000}' --feedback
```

A goal fences both the current ingress sequence and its ROS-clock admission
stamp. Only observations stamped strictly after admission may count as
feedback, even if a pre-goal DDS message is delivered after acceptance.
An uninitialized ROS clock rejects new goals; an observed backwards ROS-clock
jump aborts the active goal with `clock_reset`. Deadlines still use the
monotonic clock. Cached observations cannot produce feedback. The server admits only unit-length, finite directions in
its configured frame with advancing scene-generation/stamp and non-regressing
source generation. Explicit valid=false advisories revoke the cache and
fence older replay. A source filter selects only that source; a blank filter
accepts any source. One goal is active per server. Cancellation stops feedback
and returns `canceled`; completion reports the number of emitted updates.
A window with no fresh observations aborts rather than fabricating tracking.

This is a **bounded observation stream**, not an autonomous tracking/motion
controller or a guarantee of persistent source identity. There is no inferred
range or 3-D position. The source must be transformed to `target_frame` by
the existing TF2 bridge. Tests cover stamp replay, generation transitions,
revocation and invalid geometry; real-array tracking accuracy and physical
motion admission remain future M3 hardware gates.

## Live ROS 2 action acceptance

The Humble CI starts `m3_track_sound.launch.py` in a separate process and
runs `audition_tests/smoke_track_sound_graph.py` on an isolated DDS domain.
The test checks single-goal admission, source filtering, no pre-goal cache
replay or late delivery of a recent pre-goal observation, strictly advancing evidence, generation regression, invalid frames,
explicit retirement and subsequent new-generation recovery. It also checks
feedback counts, timeout without fresh observations, cancellation and invalid
goal rejection. The test publishes synthetic unit bearings and does **not**
validate physical localization or command robot motion.

Run the same graph test locally after `colcon build` and sourcing the
workspace by starting the namespaced launch and executing the script with
`ROS_DOMAIN_ID=119` in both terminals.

## Strict advisory admission (M3 follow-up)

The TrackSound server rejects invalid ROS timestamps (zero, negative seconds
or nanoseconds outside the canonical [0, 1e9) range) **before** updating its
persistent watermark, including for `valid=false` retirement advisories.
This prevents malformed future-dated invalidations from suppressing later
legitimate observations. Nonempty source identities are limited to 256 UTF-8
bytes for both incoming advisories and requested action source filters;
oversized goal identities are rejected at admission rather than silently
timing out. Empty source IDs remain valid only for explicit retirement
advisories and unfiltered action requests. Unit and live ROS graph regressions
cover malformed retirement, oversized IDs and subsequent recovery.
