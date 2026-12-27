# System 1 -> System 0. Only future targets, relative to the activation boundary.
# System 0 supplies the measured position at t = 0.
float64[] times
float64[] positions
# The source feedback tick and its original ROS timestamp (nanoseconds).
uint64 request_id
uint64 observation_id
# Apply only if this many targets have already elapsed at activation.
uint64 expected_count
# Echo these two fields for diagnostics. No task identity or raw actions.
uint64 chunk_id
uint32 source_offset
