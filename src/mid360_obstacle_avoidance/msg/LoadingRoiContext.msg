# New optional workflow telemetry; never a movement command.
std_msgs/Header header
string session_id
uint64 sequence
uint64 target_version
uint32 box_index
# idle, pickup, loading, unloading, return, complete, fault
string phase
string map_id
string reference_point
bool valid
bool direct_pose false
string reason
float64[3] point18
float64[3] point20
