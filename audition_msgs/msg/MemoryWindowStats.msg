# Distinct retained event records overlapping a window. Duration is summed
# clipped observed event time, not union of time or exposure.
uint64 distinct_events
uint64 incomplete_events
uint64 observed_duration_ns
# Zero exposure means unknown; not absence of sound.
uint64 exposure_ns
uint64 completed_starts
float64 observed_rate_per_hour
uint64[<=100] evidence_ids
bool evidence_truncated
