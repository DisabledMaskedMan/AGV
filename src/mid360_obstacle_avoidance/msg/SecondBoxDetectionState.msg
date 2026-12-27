# Atomic snapshot of one completed cloud; timer publications keep this header.
std_msgs/Header header
bool valid
bool remaining_valid
string session_id
uint64 target_version
string map_id
string position_source
string motion_source
uint64 motion_sequence
float64 remaining_distance
float64 max_x
float64 uncertainty_m
uint64 timebase
uint32 max_offset_ns
float64 cloud_span_s
bool header_timebase_agree
