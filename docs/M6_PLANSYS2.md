# M6.5 optional PlanSys2 integration

Scope: translate an explicitly acknowledged historical observer-location
revisit advisory into one reserved, temporary PDDL fact
`(heard_sound_at <acoustic_class> <zone>)`. It says where a sound was
heard in retained evidence, not that a person, object or sound is now
there. No goal, action, movement, entity creation or planning decision
is performed. SOURCE, BEARING, unknown places and incompatible scope
are rejected. M6.3 change advice is not automatically converted.

## Implementation plan

1. Implement and test the typed proposal policy and bounded SQLite lease
   journal without ROS dependencies. Check exact context including
   robot/instance, live/replay mode, clock domain/epoch, map ID/revision,
   configured memory frame, model/taxonomy/class mapping and known zone.
   Writes default disabled and require explicit confirmation. Consume
   the memory server's one-shot acknowledgement, not a user-supplied
   proposal. Verify preexisting domain signature and typed instances.
2. Implement the optional ROS service and PlanSys2 4.0.0 gateway in
   `optional/audition_plansys2` (ignored by default colcon discovery).
   Use only actual DomainExpert and ProblemExpert read/add/remove
   services; no mandatory planner dependency for the base packages.
3. Test using actual Humble generated messages, real PlanSys2 and memory
   DDS, including explicit acknowledgment, ownership, expiry, restart,
   wrong context, refused source evidence and unrelated facts.

## Ownership, clocks and failure handling

The planner must reserve `heard_sound_at(acoustic_class, zone)` for
this *single* bridge. ProblemExpert facts are a set with no per-fact
ownership/lease metadata; a competing writer cannot be safely
distinguished. Do not use this adapter with a whole-problem aggregator
that independently replaces the same predicate. Configuration binds the
private journal to the exact planner namespace/domain/predicate. Keep
that binding and use the same journal on restart. A preexisting equal
fact not created by this journal is never removed.

Store intent before any mutating RPC in a bounded owner-only SQLite
journal; acknowledged add becomes an active lease. Expiry is bounded
by the accepted proposal's context-clock deadline and by a new,
explicitly configured local monotonic advisory lease after acceptance.
The original memory server's private monotonic deadline is not
transferable; the one-shot server checks it at acceptance. A new lease
does not assert continuing acoustic evidence. Both clocks are checked,
and rollback or restart revokes active facts. Retraction is best effort
through the actual RPC; it cannot promise precise time guarantees while
the planner is unreachable. Neither expiration nor a failed RPC is an
authorization to drive.

Unknown add/remove outcomes are durable tombstones, never blindly
retried or discarded. A present fact after uncertain add is removable
only under the exclusive-writer contract and prior absent check; an
absent fact does not prove an in-flight add will never arrive. An
uncertain removal blocks re-add of the same fact until its late reply
and resulting absence are verified, or an operator stops/reinitializes
the isolated planner and resolves the journal. Restart does not
reassert old advice. Explicitly rejected adds do not establish
ownership. Read-only default makes no mutations or acceptance calls.

## Build and run the optional fixture

Normal repository builds skip the optional package via COLCON_IGNORE.
Use a separate workspace. The tested interface reference is
[PlanSys2 4.0.0 source](https://github.com/PlanSys2/ros2_planning_system/tree/7f24dc1420e7e13019875196fca38a89e0c6a44f)
and [released Humble messages](https://github.com/ros2-gbp/ros2_planning_system-release/tree/6675721a1c79f91b2bc37300247c57a4e153c37d).
The domain predicate listing returns names only in this release;
the adapter separately queries GetNodeDetails for exact formal types.
See the optional CI for signed apt dependencies and pinned versions.

```sh
# From an installed ROS 2 Humble environment with the optional dependencies.
mkdir -p /tmp/advisory_ws/src
cp -a audition_msgs audition_memory optional/audition_plansys2 /tmp/advisory_ws/src/
rm /tmp/advisory_ws/src/audition_plansys2/COLCON_IGNORE
(cd /tmp/advisory_ws && colcon build --packages-up-to audition_plansys2 audition_memory)
source /tmp/advisory_ws/install/setup.bash
# Run in an isolated DDS domain; actual memory, TF and PlanSys2 fixtures.
ROS_DOMAIN_ID=118 python3 optional/audition_plansys2/test/smoke_plansys2.py
```

For a custom deployment, reserve the exact predicate and instances,
configure an explicit YAML mapping and matching memory context,
and create an owner-only directory for the journal (e.g. `mkdir -m 700`).
The node starts read-only unless `enable_writes:=true` is provided.
The fixture config uses a replay simulation clock; a live config must
use the actual matching memory context and ROS clock.

```sh
ros2 run audition_plansys2 plansys2_node --ros-args -r __ns:=/advisory \
  -p config_path:=/absolute/advisory.yaml \
  -p journal_path:=/private/advisory/leases.sqlite
# Inspect durable reconciliation status.
ros2 service call /advisory/memory_plansys2/status std_srvs/srv/Trigger '{}'
# The apply service also requires the configured exact context, proposal ID
# returned by the running memory/revisit_proposals service, and confirm_write.
ros2 interface show audition_plansys2/srv/ApplyMemoryRevisitFact
```

No unauthenticated ROS request can be treated as operator identity.
Enable this only on an appropriately controlled ROS graph; the Boolean
confirmation is an explicit application boundary, not authentication.
Status reports unresolved tombstones and conflicts; they block further
new facts rather than being hidden. A startup in read-only mode never
mutates an old journal's owned facts: use the original exclusive
planner binding with writes enabled to reconcile. A planner outage
or abrupt node stop can leave a fact until cleanup is possible.
No exact external TTL or safety guarantee is claimed. The lease table
is bounded to 64 entries and reconciliation sweeps handle at most four
entries fairly per tick; RPC waits are bounded.

**Acceptance status: SOFTWARE PASS** at `8e6608dca3db572f66f4960184aee699d3ee7135`.
[Optional Humble CI 52519196712](https://github.com/ARDev1161/audition_ros2/actions/runs/52519196712)
verified exact PlanSys2 4.0.0 package installation, base discovery without
the adapter, 48 build/test results with zero errors/failures/skips and
the real DDS/PlanSys2 graph including dual-clock expiry, restart and
ownership. Both standard Humble CI runs and all three native integration
workflows passed. No physical robot/field acceptance or motion claim.
