# Optional independent provider input. Exact context and source/event identity
# required; diagnostic candidates are never consumed through this interface.
# Location is BEARING (unit direction + origin in its original frame) or
# SOURCE (position in configured map frame + finite PSD covariance).
string robot_id
string instance
string mode
string clock_domain
string clock_epoch
string map_id
string map_revision
string scene_session_id
string event_id
string source_id
uint64 source_generation
MemoryLocation location
