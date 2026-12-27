# Header copied from /robot/observation, including its frame and capture time.
std_msgs/Header header
# In this demo the observation ID is its original stamp in nanoseconds.
uint64 observation_id
uint64 chunk_id
builtin_interfaces/Time generated_at
# Relative displacements in execution order.
uint32 MAX_ACTIONS=50
geometry_msgs/Vector3[<=50] actions
# Snapshot taken by Robot, followed by local monotonic inference timings.
uint64 execution_epoch
uint64 request_id
uint64 observed_count
float64 observed_position
uint64 captured_monotonic_ns
uint64 inference_start_ns
uint64 inference_end_ns
