# Historical advisory only; no motion authorization or current-source claim.
string proposal_id
string robot_id
string instance
string mode
string clock_domain
string clock_epoch
string map_id
string map_revision
string class_label
string taxonomy_version
string model_id
# OBSERVER is where the event was heard; SOURCE is separately verified.
MemoryLocation location
uint64[<=100] evidence_ids
string reason
int64 oldest_observed_start_ns
int64 latest_observed_start_ns
int64 issued_context_ns
int64 expires_context_ns
# Also bounded by a server-local monotonic deadline, not transferable.
uint32 ttl_ms
