# Receipt freshness is separate from unverified controller SLAM sample freshness.
std_msgs/Header header
string source_id
uint64 sequence
string map_id
string reference_point
float64 x
float64 y
float64 yaw
bool valid
bool binding_invalidated
string reason
int32 localization_state
float64 acquisition_seconds
