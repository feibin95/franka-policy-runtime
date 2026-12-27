# Integrated Robot emits a snapshot every physics tick; counts refer to due waypoints.
uint64 request_id
uint64 observation_id
uint64 chunk_id
uint32 executed_count
uint32 action_count
uint64 total_executed_count
uint32 source_index
float64 position
builtin_interfaces/Time timestamp
uint64 executed_monotonic_ns
# End-of-step state and reference. Force was applied over the preceding interval.
uint64 control_tick
# First active control tick after start/reset, zero while holding.
uint64 motion_start_tick
float64 trajectory_time_s
uint32 remaining_count
float64 remaining_time_s
bool waiting_for_chunk
float64 reference_position
float64 reference_velocity
float64 velocity
float64 position_error
float64 velocity_error
float64 force
