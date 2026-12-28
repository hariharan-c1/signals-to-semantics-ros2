uint8 CLOSURE_READY=0
uint8 CLOSURE_CAPACITY_LIMIT=1
uint8 CLOSURE_END_OF_INPUT=2

std_msgs/Header header
uint64 window_id
BrakeEvent event
builtin_interfaces/Time requested_start_time
builtin_interfaces/Time requested_end_time
uint8 closure
bool complete
bool start_covered
bool end_covered
bool gap_observed
bool truncated
int64 max_input_gap_ns
EgoState[] ego_states
