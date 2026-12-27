# Same observation header and IDs as the parent ActionChunk.
std_msgs/Header header
uint64 observation_id
uint64 chunk_id
# Zero-based index into the selected window.
uint32 action_index
# Number of steps selected for dispatch, shared by all steps in this round.
uint32 action_count
geometry_msgs/Vector3 vector
uint64 execution_epoch
uint64 request_id
# Index into the original prediction before alignment.
uint32 source_index
